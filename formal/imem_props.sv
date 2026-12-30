// proto_imem: a word that was written is read, whatever was written elsewhere, until it is written again.  core_env.sv replaces the store by any words at all, so the proofs of the
// threads do not need this; but that a thread executes what the host has loaded does.
// One address, any, is followed.  It is every address at once, because the solver chooses.
`default_nettype none
`include "sva.svh"

module imem_props #(
    parameter int AW = 6
) (
    input wire          clk, we,
    input wire [AW-1:0] waddr, raddr,
    input wire [31:0]   wdata, rdata,
    input wire [31:0]   mem [0:(1<<AW)-1]
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = 1'b1;                                               // not `started`: `live` alone says that there was a write

    logic          pick, live = 1'b0;
    any_value u_pick (.Y(pick));
    logic [AW-1:0] a;
    logic [31:0]   word;
    always_ff @(posedge clk)
        if (we && pick && !live) {live, a, word} <= {1'b1, waddr, wdata};
        else if (we && live && waddr == a) word <= wdata;
    `IF_THEN(a_mem, live, mem[a] == word)
    `IF_NEXT(a_read, live && raddr == a, rdata == $past(word))       // one clock later, and if it is written in the same clock, the word from before
    `IF_NEXT(a_same, 1'b1, rdata == $past(mem[raddr]))
    `REACH(c_both, live && we && waddr == a && raddr == a && wdata != word)
    `REACH(c_other, $past(live && we && waddr != a) && live && raddr == a)
endmodule

bind proto_imem imem_props #(.AW(AW)) u_imem_props (.*);

`default_nettype wire
