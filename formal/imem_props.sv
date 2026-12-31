// proto_imem with IHP's model of its SRAM macros: a word that was written is read, whatever was written elsewhere, until it is written again.  core_env.sv replaces
// the store by any words at all, so the proofs of the threads do not need this; but that a thread executes what the host has loaded does.
// One address, any, is followed.  It is every address at once, because the solver chooses.
`default_nettype none
`include "sva.svh"

module imem_props #(
    parameter int AW = 6
) (
    input wire          clk, we,
    input wire [AW-1:0] addr,
    input wire [31:0]   wdata, rdata,
    input wire [15:0]   hi [0:63], lo [0:63],
    input wire [1:0]    dly
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = 1'b1;                                               // not `started`: `live` alone says that there was a write

    logic          pick, live = 1'b0;
    any_value u_pick (.Y(pick));
    logic [AW-1:0] a;
    logic [31:0]   word;
    always_ff @(posedge clk)
        if (we && pick && !live) {live, a, word} <= {1'b1, addr, wdata};
        else if (we && live && addr == a) word <= wdata;
    wire  [31:0]   held = {hi[a], lo[a]};
    `IF_THEN(a_mem, live, held == word)
    `IF_NEXT(a_read, live && !we && addr == a, rdata == $past(word))
    `IF_NEXT(a_keep, started && we, rdata == $past(rdata))          // a write leaves the output as it is
    `ALWAYS(a_dly, dly == 2'b11)                                    // the datasheet allows nothing else, and no function of the model depends on it
    `REACH(c_other, $past(live && we && addr != a) && live && !we && addr == a)
    `REACH(c_again, live && we && addr == a && wdata != word)
endmodule

bind proto_imem imem_props #(.AW(AW)) u_imem_props (.hi(u_hi.i_SRAM_1P_behavioral.memory), .lo(u_lo.i_SRAM_1P_behavioral.memory), .dly({u_hi.A_DLY, u_lo.A_DLY}), .*);

`default_nettype wire
