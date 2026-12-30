// proto_fifo: first in, first out, nothing lost, nothing invented.  Bound to every instance, so proto_core proves it for its four FIFOs as well.
// Every input is free in every clock, also the reset.  All of it is inductive: it holds for ever, not for a number of clocks.
`default_nettype none
`include "sva.svh"

module fifo_props #(
    parameter int W  = 8,
    parameter int AW = 3
) (
    input wire          clk, rst_n, wr_en, rd_en, empty, full,
    input wire  [W-1:0] wr_data, rd_data,
    input wire  [AW:0]  count, wp, rp,
    input wire  [W-1:0] mem [0:(1<<AW)-1]
);
    localparam logic [AW:0] DEPTH = (AW+1)'(1 << AW);

    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;
    always_comb if (!started) assume (!rst_n);

    // what docs/ISA.md says: a write into a full FIFO is dropped, even if a byte is read in the same clock; a read of an empty one does nothing
    logic [AW:0] level;
    wire wr = wr_en && level != DEPTH;
    wire rd = rd_en && level != '0;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) level <= '0;
        else        level <= level + (AW+1)'(wr) - (AW+1)'(rd);

    `ALWAYS(a_count, count == level && level <= DEPTH)
    `ALWAYS(a_empty, empty == (level == '0))
    `ALWAYS(a_full, full == (level == DEPTH))

    // One write, any one, is followed on its way through: `ahead` words have to leave before it.  It is every word at once, because the solver chooses.
    logic pick;
    any_value u_pick (.Y(pick));
    logic         live;
    logic [W-1:0] val;
    logic [AW:0]  ahead;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            live  <= 1'b0;
            val   <= '0;
            ahead <= '0;
        end else if (!live) begin
            if (wr && pick) begin
                live  <= 1'b1;
                val   <= wr_data;
                ahead <= level - (AW+1)'(rd);
            end
        end else if (rd) begin
            if (ahead == '0) live <= 1'b0;
            else             ahead <= ahead - 1'b1;
        end

    wire [AW-1:0] slot = rp[AW-1:0] + ahead[AW-1:0];
    `IF_THEN(a_order, live && ahead == '0, !empty && rd_data == val)
    `IF_THEN(a_kept, live, ahead < level && mem[slot] == val)     // makes a_order inductive

    `IF_NEXT(a_head, level != '0 && !rd, !empty && rd_data == $past(rd_data))                 // the oldest byte stays until it is read: host_props.sv needs it

    // a scenario for each corner: without them a wrong assumption could make everything above true
    `REACH(c_full, full && rd_en)
`ifdef FIFO_ALONE                           // in proto_core a thread never writes into a full FIFO: handshake_props.sv
    `REACH(c_refuse, full && wr_en && rd_en)
`endif
    `REACH(c_wrap, live && ahead == '0 && rd && wp[AW] && rp[AW])
    `REACH(c_last, live && ahead == DEPTH - 1'b1)
    `REACH(c_again, empty && wp == DEPTH)
endmodule

bind proto_fifo fifo_props #(.W(W), .AW(AW)) u_fifo_props (.*);

`default_nettype wire
