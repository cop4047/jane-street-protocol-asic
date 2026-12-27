// First-word-fall-through FIFO for one clock, adapted from mdp_fifo of the fpga-pipeline library.
// The rules are the same: a write while full is dropped even if a word is read in the same clock, a read while empty does nothing.
// The head register of the FPGA version is gone: eight words are an 8:1 multiplexer here, not a RAM.
`default_nettype none

module proto_fifo #(
    parameter int W  = 8,
    parameter int AW = 3
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          wr_en,
    input  wire  [W-1:0] wr_data,
    input  wire          rd_en,
    output logic [W-1:0] rd_data,      // valid while !empty
    output logic         empty,
    output logic         full,
    output logic [AW:0]  count
);
    logic [W-1:0] mem [0:(1<<AW)-1];
    logic [AW:0]  wp, rp;

    assign count   = wp - rp;
    assign empty   = (wp == rp);
    assign full    = (wp == {~rp[AW], rp[AW-1:0]});
    assign rd_data = mem[rp[AW-1:0]];

    always_ff @(posedge clk)
        if (wr_en && !full) mem[wp[AW-1:0]] <= wr_data;

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            wp <= '0;
            rp <= '0;
        end else begin
            if (wr_en && !full)  wp <= wp + 1'b1;
            if (rd_en && !empty) rp <= rp + 1'b1;
        end
endmodule

`default_nettype wire
